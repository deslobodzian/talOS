# Autonomous (`frc/autonomous`)

Zero-allocation (`REQ-RT-06`) building blocks for FRC autonomous routines:
[action.h](action.h) (`AutoAction`, `ActionRegistry`),
[routine_runner.h](routine_runner.h) (`RoutineRunner`),
[field_mirror.h](field_mirror.h), [selection.h](selection.h), and
[progress.h](progress.h).

## Quick start: register C++ actions and run Studio Auto routines

Register actions once in your autonomous node's constructor (never inside
`update()`), compile routines against your loaded paths/trajectories/poses,
and step `RoutineRunner` each tick:

```cpp
#include "frc/autonomous/action.h"
#include "frc/autonomous/routine_runner.h"

// 1. Register custom C++ actions at startup (subclass AutoAction for complex
//    state machines, or use RegisterFn / RegisterInstant for concise hooks).
frc::autonomous::ActionRegistry actions;
actions.RegisterFn(
    "intake_collect", "Run intake roller until sensor detects a piece",
    [&](const frc::autonomous::ActionContext&) { intake_lane.send(kIntakeTarget); },
    [&](const frc::autonomous::ActionContext&) {
      intake_lane.send(kIntakeTarget);
      return intake_state->has_piece()
                 ? frc::autonomous::ActionStatus::kSucceeded
                 : frc::autonomous::ActionStatus::kRunning;
    },
    [&](const frc::autonomous::ActionContext&) { intake_lane.release(); },
    /*subsystem=*/"intake", /*default_timeout_s=*/2.0);

actions.RegisterInstant(
    "release_piece", "Release piece from manipulator",
    [&] { manipulator_lane.send(kReleaseTarget); }, /*subsystem=*/"manipulator");

// Optional: export auto_actions.json for Studio Auto autocomplete.
const std::string manifest_json = actions.ExportManifestJson();

// 2. Compile routines once at startup (fails closed on missing assets/actions).
frc::autonomous::RoutineAssets assets;
assets.paths["to_pickup"] = loaded_spatial_path;  // from .path.json
assets.poses["score_pose"] = blue_score_pose;
assets.field_mirror = frc::autonomous::FieldMirror{field_config};
assets.actions = &actions;

std::string error;
auto runner = frc::autonomous::RoutineRunner::Create(specs, assets, cfg, &error);
if (!runner) {
  throw std::runtime_error(error);  // fail closed before the match
}

// 3. On autonomous start (latches `is_red_alliance` for the entire routine
//    run) and each update() tick (zero heap allocations):
runner->Start(selected_index, node.monotonic_now(), is_red_alliance);
const auto out = runner->Step({
    .now = node.monotonic_now(),
    .pose = estimated_pose,
    .vx_mps = drive_state->vx_mps(),
    .vy_mps = drive_state->vy_mps(),
    .omega_radps = drive_state->omega_radps(),
    .pose_valid = pose_is_valid,
});
if (out.drive.active) {
  chassis_lane.send(drivetrain::ChassisTarget{
      out.drive.vx_mps, out.drive.vy_mps, out.drive.omega_radps});
}
```

## Calling your actions from Studio Auto (`autonomous.toml` & `.path.json`)

Every registered action name is directly callable from routine steps
([routine_grammar.h](../trajectory/routine_grammar.h)) and spatial path event
markers:

```toml
[subsystem.routine.two_piece]
steps = [
  "start intake_collect",
  "mpcc to_pickup",
  "deadline drive_to score_pose & do intake_collect timeout 1.5",
  "do release_piece",
  "stop intake_collect",
]
```

Inside a `.path.json` event marker's `"action"` field, use a bare action name
(`"intake_collect"`, equivalent to `start intake_collect`) or an explicit
`start <action>`, `do <action> [timeout <s>]`, or `stop <target>` step.

## Safety and real-time contracts

- **Fail-closed compilation:** Unknown paths, trajectories, split indices,
  poses, actions (including inside `.path.json` event markers), and dual-motion
  compound steps are rejected by `RoutineRunner::Compile()`.
- **Zero per-tick allocation (`REQ-RT-06`):** Splits, red-alliance flips, and
  straight-line trajectory storage are pre-allocated at startup; `Start()`,
  `Step()`, `Cancel()`, and `Reset()` allocate nothing.
- **Latched alliance per run:** `Start(routine_index, now, alliance_red)`
  latches the alliance for the entire routine run (driving pre-flipped paths,
  trajectories, poses, and `ActionContext::alliance_red` on every tick).
- **Neutral on lost pose:** When `pose_valid` is `false` (or kinematics are
  non-finite) during a motion step, `Step()` outputs `drive.active = false`
  without advancing the motion step.
