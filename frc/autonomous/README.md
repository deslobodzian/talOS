# Autonomous (`frc/autonomous`)

Zero-allocation (`REQ-RT-06`) building blocks for FRC autonomous routines:
[auto_coordinator.h](auto_coordinator.h) (`AutoCoordinator`),
[drive_controller.h](drive_controller.h) (`DriveController`),
[match_session.h](match_session.h) (`MatchSession`, `ActiveTimer`, `MatchProgress`),
[params.h](params.h) (validated parameter & motor-limit helpers),
[action.h](action.h) (`AutoAction`, `ActionRegistry`),
[routine_runner.h](routine_runner.h) (`RoutineRunner`),
[field_mirror.h](field_mirror.h), [selection.h](selection.h), and
[progress.h](progress.h).

## Quick start: compose `AutoCoordinator` in a robot node

`AutoCoordinator` is a library component (like `SwerveDrivetrain` and
`TeleopDrive`): it owns no topics, `TargetLane`s, or `DriverStation` handles.
Your robot node owns its subscriptions, lanes, and state publishers, passes
`ds`, `pose`, and `now` into `Step()`, and flushes lanes only when
`result.active` is `true`:

```cpp
#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "frc/autonomous/auto_coordinator.h"
#include "frc/autonomous/params.h"

class Autonomous {
 public:
  explicit Autonomous(talos::Node& node)
      : node_{node},
        pose_{node.subscribe<geometry::PoseEstimate>("/pose_estimator/state")},
        drive_{node, "drivetrain", "auto"},
        ds_{node},
        state_{node.publish<autonomous::AutonomousState>(autonomous::topics::kState)},
        status_{node.publish<autonomous::AutonomousStatus>(autonomous::topics::kStatus)},
        coordinator_{node, MakeOptions()} {}

  void update() {
    const auto res = coordinator_.Step(ds_, pose_, node_.now());
    if (res.active && res.drive.active) {
      drive_.send(drivetrain::ChassisTarget{
          res.drive.vx_mps, res.drive.vy_mps, res.drive.omega_radps});
    } else {
      drive_.release();
    }
    state_.send(autonomous::AutonomousState{
        res.phase, res.routine_index, res.step_index});
    status_.send(autonomous::AutonomousStatus{res.start_pose_mismatch});
  }
};
```

## Registering C++ actions and running Studio Auto routines

Register actions inside `AutoCoordinatorOptions::register_actions` (or directly
on an `ActionRegistry` when driving `RoutineRunner` standalone), compile
routines once at startup, and step each tick with zero heap allocations:

```cpp
#include "frc/autonomous/action.h"
#include "frc/autonomous/routine_runner.h"

frc::autonomous::ActionRegistry actions;
actions.RegisterFn(
    "collect_piece", "Run mechanism until piece sensor detects a piece",
    [&](const frc::autonomous::ActionContext&) { stage_collect(); },
    [&](const frc::autonomous::ActionContext&) {
      stage_collect();
      return sensor_has_piece()
                 ? frc::autonomous::ActionStatus::kSucceeded
                 : frc::autonomous::ActionStatus::kRunning;
    },
    [&](const frc::autonomous::ActionContext&) { release_mechanism(); },
    /*subsystem=*/"collector", /*default_timeout_s=*/2.0);

actions.RegisterInstant(
    "release_piece", "Release piece from manipulator",
    [&] { stage_release(); }, /*subsystem=*/"manipulator");

// Optional: export auto_actions.json for Studio Auto autocomplete.
const std::string manifest_json = actions.ExportManifestJson();
```

## Field frame

Poses, paths and gates use WPILib's centre-origin field frame: origin at the field
centre, +X toward the Blue alliance wall, +Y left when facing +X, yaw
counter-clockwise. A robot facing away from the Blue wall has yaw π.

`.path.json` files in this frame are `"version": 2`. Version 1 files measured
from the Blue corner and are refused; convert each one once with
`python3 tools/convert_path_to_field_centre.py --help`. Choreo `.traj` files
still measure from the Blue corner, and the loader converts them.

## Calling your actions from Studio Auto (`autonomous.toml` & `.path.json`)

Every registered action name is directly callable from routine steps
([routine_grammar.h](../trajectory/routine_grammar.h)) and spatial path event
markers:

```toml
[subsystem.routine.two_piece]
steps = [
  "start collect_piece",
  "mpcc to_pickup",
  "deadline drive_to score_pose & do collect_piece timeout 1.5",
  "do release_piece",
  "stop collect_piece",
]
```

A pose may set `max_linear_mps` to have `drive_to` approach it more slowly than
the routine's own limit, e.g. onto a game piece, and `position_tolerance_m` to
have it come closer than the routine's own tolerance before the step ends, e.g.
where it scores.

Inside a `.path.json` event marker's `"action"` field, use a bare action name
(`"collect_piece"`, equivalent to `start collect_piece`) or an explicit
`start <action>`, `do <action> [timeout <s>]`, or `stop <target>` step.

## Safety and real-time contracts

- **Fail-closed startup (`REQ-CONTRACT-18`):** Unknown routines, out-of-box
  poses, bad numeric parameters, missing motor limits, and uncompilable routine
  steps throw `std::invalid_argument` naming the exact key at construction.
- **Zero per-tick allocation (`REQ-RT-06`):** `AutoCoordinator::Step()`,
  `MatchSession::Persist()`, `RoutineRunner::Start()`/`Step()`/`Cancel()`/
  `Reset()`, and `Selection::get()`/`set()` allocate nothing on the loop thread.
- **Write-ahead restart safety (`REQ-SAFE-31`):** `AutoCoordinator` starts
  `INHIBITED`, persists `MatchProgress` before returning `active = true`,
  resumes an in-progress same-match routine without refiring, and holds
  `HOLD` on corrupt or signature-mismatched records until a new match.
- **Latched alliance & double-fault pose guard:** `DriveController` enforces a
  `command_timeout + 2 * period` sample-freshness bound and field usable-box
  checks; `AutoCoordinator` gates arming on configured start-pose tolerances
  and outputs `drive.active = false` whenever pose becomes unusable.
