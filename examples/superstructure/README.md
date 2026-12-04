# Superstructure example

An intake, an elevator, and a superstructure that sequences them, written as
three **separate nodes** that talk only over topics. Goals travel on target
lanes; see [target policy and safety](../../ARCHITECTURE.md).

```
 /superstructure/target/teleop ─┐
 /superstructure/target/auto   ─┴▶ superstructure ──▶ /intake/target/superstructure   ──▶ intake   (roller + beam break)
                                       ▲  ▲        ──▶ /elevator/target/superstructure ──▶ elevator (motion-magic TalonFX + bottom switch)
                                       │  └──────────── /intake/state   ◀─────────────────┘     │
                                       └─────────────── /elevator/state ◀──────────────────────┘
```

Which lanes count in which mode is config. The superstructure uses the default
`[robot.targets]` policy; the intake and elevator each replace it with a
`[targets]` table in their subsystem file, so only the superstructure drives
them, in both modes:

| Subsystem | teleop | autonomous | Set in |
|---|---|---|---|
| superstructure | `/superstructure/target/teleop` | `/superstructure/target/auto` | default `[robot.targets]` |
| intake | `/intake/target/superstructure` | `/intake/target/superstructure` | `[targets]` in `subsystems/intake.toml` |
| elevator | `/elevator/target/superstructure` | `/elevator/target/superstructure` | `[targets]` in `subsystems/elevator.toml` |


The intake and elevator are thin wrappers over
[`talOS/mechanisms`](../../talOS/mechanisms/README.md) building blocks: the
intake's roller is a `RollerWithSensor` and the elevator's lift a
`PositionMechanism`. Each node maps its own goal message to the block's
`set_goal()` (or `stop()` without a live target), calls its `update()`, and
maps the block's phase to its own status enum.

- **intake**: IDLE → INTAKING (roller in) → HOLDING once the beam breaks (small
  hold voltage) → EJECTING (reverse for `eject_us`, a required key; this
  config sets 500000 µs) → IDLE. Roller voltages are `intake_v`, `hold_v`,
  and `eject_v`, in the `[roller]` table with `sensor = "beam_break"`. An EJECT asked while IDLE
  does nothing (`idle_runs` is off). With no target (stale, released or
  never sent) it behaves as asked for IDLE with the roller neutral; the state
  machine still tracks the beam break and finishes a timed eject. Losing
  enable cancels an eject or intake in progress (back to IDLE); a held piece
  stays HOLDING. `/intake/state` (`demo.IntakeStatus`) carries `sensor_connected`
  from the beam break's `connected()` validity: while the sample is invalid,
  `sensor_connected` is false, `has_piece` keeps its last valid value, and
  INTAKING leaves the roller neutral rather than blocking indefinitely
  ([RollerWithSensor](../../talOS/mechanisms/README.md#rollerwithsensor)).
- **elevator**: motion magic to the goal height (clamped to
  `min_rot`..`max_rot`, 0..12, in the `[lift]` table) while it has a target. It reports STOWED at 0, MOVING,
  or AT_GOAL (within `tolerance_rot`), and echoes the goal that `at_goal`
  refers to. With no target the lift is neutral (it never holds an old goal);
  its status echoes goal 0 with `at_goal` false, and reads STOWED within
  `tolerance_rot` of 0, MOVING elsewhere. See [Homing](#homing) for HOMING and
  HOMING_FAILED. A goal above `max_rot` is clamped and echoed as
  `max_rot`, so a `high_rot` set above it keeps the superstructure in
  RAISING, waiting for a height it never asked for.
- **superstructure**: STOWED → INTAKING (on INTAKE) → HOLDING (the intake
  has the piece) → RAISING (on SCORE_HIGH, elevator to `high_rot`) → SCORING
  (the elevator is at that height; intake ejects) → STOWED (the piece is gone).
  Cancellation is checked every tick: STOW or no goal (disabled, stale, released
  or never sent) abandons the active sequence immediately. With fresh mechanism
  statuses it requests intake IDLE and elevator height 0. If either status is
  stale, it releases **both** mechanism lanes instead of renewing a high
  elevator goal or EJECT. The mechanisms then have no target and are neutral;
  this is not a gravity-compensating elevator hold. The reported sequence falls
  back to HOLDING only when a fresh intake status with `sensor_connected` still
  sees a piece, otherwise STOWED; a disconnected beam break does not hold or
  score on `RollerWithSensor`'s latched `has_piece`. Once both statuses return,
  sequencing starts from those observations
  and the current command, not the interrupted step: a piece that left during
  the outage is not scored again. Normal sequencing republishes both lanes
  every tick.

Every tunable (voltages, eject time, tolerance, heights, homing) is a parameter read
from the robot config: the intake's and elevator's by their building block
from its `[roller]` or `[lift]` table (`node.param<T>("lift.tolerance_rot")`),
the superstructure's with `node.param<T>("key")` in C++, `node.param("key")`
in Python.

The nodes are implemented once in C++ (`cpp/`) and wrapped in Python (`py/`)
via `TALOS_EXPORT_NODE` and `talos.cpp_node`, so both sets of binaries and
tests run the exact same implementation without duplicating logic.

For node APIs and message/build conventions, see the
[node development guide](../../docs/NODE_DEVELOPMENT_GUIDE.md).

## Homing

A TalonFX counts rotations from where it powered on, and a reset (brownout,
CAN fault) restarts that count at 0 wherever the carriage is. A goal of 10 in
that frame is 10 rotations above the carriage, not 10 above the bottom. So
heights count from a bottom limit switch (`[digital_inputs.bottom_limit]`,
named by `[lift] limit_switch` with `homing = "limit_switch"`), and the lift keeps the default `position_frame = "rezero"`: the devices layer
sends its motion-magic goals neutral until `Motor::rezero` has zeroed it, and
again whenever a TalonFX reset or a RoboRIO reboot drops that zero
(`zeroed()` false; see the node development guide's rezero paragraph).

The switch is normally open and wired between the DIO signal pin and ground.
The RoboRIO input's pull-up reads true while the carriage is off it and false
once the carriage closes it, so the elevator takes "at the bottom" from a
false reading. A cut or unplugged wire then reads "not at the bottom": homing
fails instead of zeroing the lift mid-travel and then driving it past the top.

While unzeroed the elevator reports HOMING, with `goal_rot` 0 and `at_goal`
false. With a live, finite target it drives the lift down at `homing_v` volts
(negative: down, toward the switch), a voltage request, which a dropped zero
does not hold and which the TalonFX bounds by the lift's current and voltage
limits. Once the switch has read closed on `home_samples` consecutive elevator
periods (default 3) it calls `rezero(0)`; until then homing keeps driving,
and any open reading, or a sample that is not `connected()`, restarts the
count, so a one-tick glitch mid-travel does not zero the lift partway up.
It goes on to the target's goal in the same tick only if the lift is already
at rest (slower than `homing_stall_rps` on its last `home_samples` velocity
samples); otherwise it stays HOMING, neutral, until it is, so the first
motion-magic move starts from rest instead of from the homing speed, which
would carry the lift past the switch
([settling](../../talOS/mechanisms/README.md#positionmechanism)).
A lift already resting on the switch zeroes there without moving, whether or
not the robot is enabled.

HOMING_FAILED latches, neutral, in three cases:

- the switch has not closed within `homing_timeout_us` of the first homing
  command (time with no target counts too), or the zeroed lift has not come
  to rest within `homing_timeout_us` of the first target after the zero;
- the lift has moved slower than `homing_stall_rps` for `homing_stall_us`
  while homing pushes it (jammed, or the motor is not turning);
- the switch reads closed while the zeroed lift is more than
  `home_margin_rot` above 0 (stuck closed or shorted), which the first move up
  after the zero shows.

It clears only when the Driver Station reports disabled; the next enabled
target retries. A stale hardware link, which also makes `robot_enabled` false,
does not clear it. The constructor refuses a `homing_v` that does not point
down toward `home_rot` at `min_rot` (0) or exceeds half the lift's
`max_voltage`, a `max_rot` not finite or not above `min_rot`, a
`homing_timeout_us`, `homing_stall_rps`, `homing_stall_us` or
`home_margin_rot` that is not positive and finite, and a `home_samples` below
1. These are `PositionMechanism`'s limit-switch homing rules
([talOS/mechanisms](../../talOS/mechanisms/README.md#positionmechanism)).

Homing runs on any live target while unzeroed rather than on a separate
operator request. Like every other motion it needs `robot_enabled` and a
non-null `Target::get()`, so a disabled robot or a stale, released or
never-sent lane moves nothing. An unzeroed elevator cannot serve any goal, the
move is down, toward the stowed position the superstructure falls back to,
slowly and time-bounded, and a separate request would leave an autonomous
routine or a mid-match reset stuck until a driver noticed.

The lift has no hardware soft limits (`soft_limits = false`), and config
load refuses `soft_limits = true` on its `"rezero"` frame. The gateway checks
soft limits only against position and motion-magic demands and passes
duty-cycle and voltage requests, but the TalonFX (and the physics simulator)
enforces them on the measured position in every control mode, in its
power-on frame, from thresholds the RoboRIO applies once with the static
motor config; no request carries them, so no rezero moves them. After a reset
at height the reverse limit of 0 sits at the carriage, so it would stop
homing at once, and the forward limit would allow travel past the top.
`max_rot` bounds goals in the homed frame instead.

In software that clamp is the only protection at the top of travel: it bounds
the goals, not a carriage that overshoots, coasts or is driven by a bad gain.
So the lift declares `forward_limit_switch = "NormallyOpen"`: a switch wired
to the TalonFX's own forward limit input stops upward output in every control
mode, whatever the frame (see [talOS/hardware](../../talOS/hardware/README.md)).
That is also Phoenix's default, so with no switch wired nothing changes; use
`"NormallyClosed"` for a switch that also stops the lift when its wire breaks.

## Layout

```
messages/          shared by the C++ and Python nodes
  intake.fbs  elevator.fbs  superstructure.fbs   namespace demo; structs + enums
  BUILD                                          talos_messages(topics = {...}, include_prefix = "demo")
config/
  subsystems/      intake.toml  elevator.toml  superstructure.toml: devices + params;
                   telemetry.toml: the telemetry node's subsystem
  robot.toml       the example robot's manifest, launching cpp/
  robot_py.toml    the same manifest, launching py/ (only the `node =` lines differ)
cpp/               the C++ node implementations, shared library, and test
py/                Python wrappers (via talos.cpp_node) and Python Sim test
```

## Test it

```sh
bazel test //examples/superstructure/...
```

`cpp/superstructure_test.cc` runs all three nodes in one `talos::testing::Sim`,
with `SimHardware` standing in for the bridge and the Driver Station (enabled,
in teleop) and `config/robot.toml` as the config. It walks the whole sequence
by publishing the driver's goal on `/superstructure/target/teleop`
(`PublishTarget`) and flipping the beam break, and it checks the roller
voltages, the elevator's motion-magic demand, `at_goal`, the eject, and the
return to STOWED. It also checks that disabling the robot neutralizes every
motor (the superstructure, losing its own goal, steps back to HOLDING), that a
missing, released or stale goal counts as STOW, and that stale mechanism
statuses release both lanes. Coordinator-only tests cover STOW during stale
RAISING, EJECT release during SCORING when either dependency goes stale,
release/disable/goal expiry with stale statuses, and recovery from fresh
observations without replaying a completed score, and the superstructure
alone also ignores a lane of a source its `[targets]` does not list and a
goal of an earlier Driver Station generation, refuses a bad `high_rot`, and
allocates nothing per tick. The elevator carries every case of the node test
matrix ([TESTING.md §7](../../docs/TESTING.md#7-the-node-test-matrix)):
it goes neutral on a stale, released or never-sent lane, while disabled, on
Driver Station loss, with the lift disconnected, on a non-finite goal, on a
live lane of a source its `[targets]` does not list and on a goal stamped
with an earlier Driver Station generation, allocates nothing per tick, and
clamps goals to its travel at both ends. Its homing tests start it unzeroed
and home it on a live target before it reaches the goal, keep homing through a
one-tick closed reading mid-travel, re-home it after
`SimHardware::reset_device` at height without applying a motion-magic goal in
the restarted frame, keep it still while disabled or with a non-finite,
stale, released or never-sent lane, and latch HOMING_FAILED on the timeout
(kept through a stale-link glitch, cleared by a Driver Station disable), on a
stall and on a switch stuck closed. Its bad-parameter case refuses unsafe
homing parameters, naming the key. The other tests start the lift on its closed
switch, which reads false. The intake carries the matrix's cases but the
disconnected-feedback and non-finite ones: it drives at a live lane, goes
neutral while disabled, on a stale lane (keeping its state), a released or
never-sent lane, Driver Station loss, a lane of a source its `[targets]`
does not list and a goal of an earlier generation, refuses a bad `[roller]`
parameter naming the key and allocates nothing per tick; for its sensor it
clears `sensor_connected` with a neutral roller when the beam break
disconnects until it reconnects, and it ejects for `eject_us` in
microseconds. All of these are in `cpp/superstructure_test.cc`, which
`tools/check_node_matrix.py` checks as one file.
`py/superstructure_test.py` hosts the C++ nodes through `talos.cpp_node`, so
the matrix asks no case of it; it covers Python host integration, disabled
operation, target loss, beam-break disconnect, a goal of an earlier
generation and a non-finite elevator goal with `talos.testing.Sim` and
`config/robot_py.toml`; the shared C++ suite owns the detailed mechanism
scenarios.

## Run it in simulation

Check the graph first. This asks every node what it publishes and subscribes
to, lints the whole graph, and exits:

```sh
bazel build //talOS/launcher //talOS/bridge:hardware_node \
  //talOS/simulation:sim_gateway //talOS/telemetry:node \
  //examples/superstructure/cpp:all //examples/superstructure/py:all
./bazel-bin/talOS/launcher/launcher --config examples/superstructure/config/robot.toml --describe-only
```

Then run it live against the lightweight sim gateway, which stands in for the
RoboRIO and moves motors straight to their demands:

```sh
./bazel-bin/talOS/launcher/launcher --config examples/superstructure/config/robot.toml \
  --sim --start-sim-gateway --duration-s 5
```

Use `--config examples/superstructure/config/robot_py.toml` in either command
to run the Python nodes instead. Both configs declare the same graph.

The gateway supplies enabled teleop Driver Station packets by default, but
nothing in this example publishes a superstructure goal. Without a goal,
the coordinator requests intake IDLE and elevator height 0 only while both
mechanism statuses are fresh; otherwise it releases both mechanism lanes.
The lightweight gateway reports every digital input false, which the
elevator reads as its bottom switch closed, so it zeroes at once where the
lift starts. Under the RoboRIO program in WPILib simulation, an input nothing
drives reads true, as an unwired pull-up does, so there the elevator homes
until its stall or timeout stop.


## Write your own mechanism

A mechanism node is a target lane, a state publisher and the control
between them. The control can be a
[`talOS/mechanisms`](../../talOS/mechanisms/README.md) class, as in
`cpp/elevator.h` and `cpp/intake.h` (the library's README has a minimal
node), or your own code driving the node's `Motor` directly: the library
is an optional helper
([the library, or your own code](../../docs/FIRST_MECHANISM.md#9-position-mechanisms-the-library-or-your-own-code)).

Give a robot repository of your own
([first mechanism](../../docs/FIRST_MECHANISM.md#2-make-your-robot-repository))
a position-controlled wrist, from that repository's root:

```sh
bazel run @talos//tools:new_subsystem -- wrist --lang cpp --type position
```

Do not scaffold into talOS's own robots (`bench/`, these examples): a
team's mechanism belongs in its robot repository. `--dry-run` inspects the changes without writing them. Use `--lang py` for a
Python implementation. Omitting `--type position` generates a velocity
mechanism, not an angle-controlled wrist. With `new_subsystem`, adding
`--raw` to `--type position` writes the wrist's homing and limits in
`wrist.h` itself instead of using the library
([writing the arm yourself](../../talOS/mechanisms/README.md#writing-the-arm-yourself));
the rest of this section describes the library version.

The generator writes `wrist/`:

```text
BUILD
wrist_message.fbs       wrist.WristTarget(position_rot), wrist.WristState,
                        wrist.WristHoming
wrist.h                 wrist::Wrist
wrist.cc                TALOS_NODE entry point
node_test.cc
testdata/robot.toml
testdata/wrist.toml
testdata/neighbor.toml  another subsystem's motor, valid while the test
                        disconnects the wrist's
```

The package's `:messages` target uses `include_prefix = "wrist"` and declares
`/wrist/state`; its node target is `:node`. `wrist::Wrist` is a thin node
over a `talos::mechanisms::PositionMechanism` named `wrist`, as the elevator
is (see [Homing](#homing)): it passes a live target to `set_goal()`, calls
`stop()` otherwise, and maps the mechanism's phase to `/wrist/state`'s
HOMING, HOMED or FAILED. The mechanism does the rest, with the elevator's
switch wiring, `home_samples` debounce, failure latches and parameter
checks: Motion Magic on the motor `wrist`, at goal within `tolerance_rot`, a
home switch, `wrist_home`, at the reverse end of travel that zeroes it,
`position_frame = "rezero"` holding its goals until then, and goals clamped
to `min_rot..max_rot`; the motor has no hardware soft limits.

The subsystem file is `subsystems/wrist.toml`: it contains
`node = "//wrist:node"`, a 20000 µs node period,
the mechanism's `[wrist]` parameter table, a TalonFX with the lowest unused
CAN id in `1..62` and a home switch with the lowest unused DIO channel in
`0..30` (a pin an MXP PWM output holds counts as used), both explicitly marked as placeholders. The rest of its homing
setup is placeholder too: `max_rot = 0.001` confines every target to within
0.001 rotations of the switch until you set the measured travel, and
`homing_v = -0.5` (with `homing_timeout_us`, generated as 3 s in the template) needs its
direction checked before the first enable. The generator appends the
subsystem name and path to `robot.toml` and regenerates that config's
manifest plus manifests of configs that include it. In simulation the robot
runs `robot_sim.toml`, the simulation-only config, which includes
`robot.toml`, which never reads it back; when `BUILD` can be updated, the
generator creates `robot_sim.toml`, `robot_sim_manifest.bzl`,
`sim_manifest_sync_test`, and `sim_graph_test` automatically, retargets
`talos_sim(name = "sim")` to `robot_sim.toml`, and `Next:` prints the block to
append to `robot_sim.toml` plus the `bazel run //:sim -- --duration-s ...`
command that runs it (falling back to printing `robot_sim.toml`, its manifest
command, and a `@talos//talOS/launcher` command only when `BUILD` cannot be
edited). The wrist moves there only with that
block: on a robot with no other binding, a teleop binding on button 3 (`position_rot = 1.0`), a
`[targets]` override for an autonomous policy with no writer, a simulated
travel (`max_rot`, `home_margin_rot`), a simulated home switch on `wrist_home` that closes just
below where the motor starts (`sim_motor`, `sim_closed_at_rot`; see
[the hardware README](../../talOS/hardware/README.md)), so homing drives to
it, and simulated `slot0` gains.
`subsystems/wrist.toml` keeps its binding commented and its gains zero, so
none of these values reaches the robot. `Next:`'s simulation command holds
button 3 from second 3 to second 6.

The Python variant puts `wrist.py` and `node_test.py` in the same package,
not in a separate `py/` directory. It uses the same schema, `:node` target
and subsystem file, and is the same thin node over
`talos.mechanisms.PositionMechanism` (`//talOS/python:mechanisms`), the
C++ mechanism through the node API.
For implementing and wiring additional behavior, use the
[node development guide](../../docs/NODE_DEVELOPMENT_GUIDE.md).


