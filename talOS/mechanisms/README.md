# talOS/mechanisms

Optional configured building blocks for the common FRC mechanisms: a
subsystem node that uses one is a thin wrapper (a target lane in, a state out,
and one library object that does the control, homing, readiness and fault
handling), and a node may instead drive its devices directly
([writing the arm yourself](#writing-the-arm-yourself)).
`new_subsystem --type position` generates a node on `PositionMechanism`;
with `--raw` it writes the homing and limits out in the node's own file
instead.

| Class | For | State message |
|---|---|---|
| `PositionMechanism` | elevator, arm, hood, wrist, turret | `control::PositionState` |
| `VelocityMechanism` | flywheel, roller, conveyor | `control::VelocityState` |
| `RollerWithSensor` | intake, indexer with a beam break | phase + `has_piece()` (no shared message) |

The layer sits between `talOS/devices` and robot code and uses only the
devices layer's public API (`Motor`, `DigitalInput`, `CANcoder`,
`DriverStation`, `robot_enabled`). The messages are `//talOS/msgs:control`.
A Python node composes the same classes through `talOS/node_api`'s C ABI as
`talos.mechanisms.PositionMechanism`, `VelocityMechanism` and
`RollerWithSensor` (`//talOS/python:mechanisms`, enums `PositionPhase`,
`PositionFault`, `VelocityPhase`, `RollerCommand`, `RollerPhase`): the same
method names, the getters as properties, `state()` returning the `control`
message. A Python robot can also host a whole C++ node built on them through
`TALOS_EXPORT_NODE` and `talos.cpp_node`, as `examples/superstructure/py/`
does.

```python
from control.PositionTarget import PositionTarget
from control.PositionState import PositionState
import talos
from talos.mechanisms import PositionMechanism

class Wrist:
    def __init__(self, node):
        self.wrist = PositionMechanism(node, "wrist")
        self.target = talos.Target(node, PositionTarget)
        self.state = node.publish(PositionState, "state")

    def update(self):
        t = self.target.get()
        if t is not None:
            self.wrist.set_goal(t.position_rot, t.feedforward_v)
        else:
            self.wrist.stop()
        self.wrist.update()
        self.state.send(self.wrist.state())
```

Build it with `talos_py_node(..., deps = ["//talOS/python:mechanisms"])`.

## Using one

Each class is a member of a node, constructed from the `talos::Node&` and a
name. The name is both the motor (`[motors.<name>]`) and the parameter table
(`[<name>]` in the subsystem file, `[subsystems.<sub>.<name>]` in a
single-file config). Every tick the node calls `set_goal(...)` (or `hold()`)
only while its `talos::Target` is live, otherwise `stop()`, then `update()`:

```cpp
#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/position_mechanism.h"

class Wrist {
 public:
  explicit Wrist(talos::Node& node)
      : wrist_{node, "wrist"},
        target_{node},
        state_{node.publish<control::PositionState>("state")} {}
  void update() {
    if (const control::PositionTarget* t = target_.get()) {
      wrist_.set_goal(t->position_rot(), t->feedforward_v());
    } else {
      wrist_.stop();
    }
    wrist_.update();
    state_.send(wrist_.state());
  }

 private:
  talos::mechanisms::PositionMechanism wrist_;
  talos::Target<control::PositionTarget> target_;
  talos::Publisher<control::PositionState> state_;
};
TALOS_NODE(Wrist)
```

```toml
[subsystem]
name = "wrist"

[wrist]
tolerance_rot = 0.01
min_rot = 0.0          # a homed mechanism needs a finite travel
max_rot = 0.4          # inside the sensor rotation around offset 0
absolute_margin_rot = 0.05  # hard stops and overshoot beyond the travel
homing = "absolute"
absolute_sensor = "angle"

[motors.wrist]
can_id = 3

[sensors.angle]
type = "CANcoder"
can_id = 4
```

Build it with `talos_cc_node(..., deps = ["//talOS/mechanisms", "//talOS/msgs:control"])`.
`examples/superstructure/cpp/elevator.h` and `intake.h` are complete nodes
built this way.

## Safety

The framework's rules hold unchanged (ARCHITECTURE.md "The tick"). A request
(`set_goal`, `hold`, `stop`, `clear_fault`) is accepted only inside the
node's `update()`; from the constructor, `every()` or a message callback it
throws `std::logic_error` naming the mechanism, as a `Motor` setter does
(`talos::RequireInUpdate`). It lasts only the tick it was made in: the
mechanism's `update()` in that same tick consumes it, and one left from a
tick whose `update()` was skipped is dropped. So a tick without `set_goal()`
drives nothing and the devices layer sends neutral. The library never
actuates on its own: no hold after the target goes, no spin-down without a
goal, no homing without a goal. It also drives nothing while
`robot_enabled(node)` is false or on a non-finite goal or feedforward;
`PositionMechanism` and `VelocityMechanism` drive nothing with a
disconnected motor, while `RollerWithSensor` reads no motor feedback and
relies on the gateway, which neutralizes a motor whose feedback is invalid.
It does not read a lane itself: gating on a live `Target` is the owner's call,
as in the example above, and the devices flush enforces it too (REQ-SAFE-41).

A node that stalls (more than two of its periods between `update()` ticks:
a stopped process, an overrunning tick) observes nothing meanwhile, and the
bridge's owner timeout may send its motors neutral. So no time of such a
gap beyond two periods counts toward what permits an action: the stall-homing
stillness, at-goal and
piece debounces count two periods of it (ticks persistently that far apart
still confirm, more slowly), and at speed starts its count over; a
stall-homing push stays active across gaps within the owner timeout and
starts over only on `HardwareLink::output_interruptions()`. What stops or faults (the homing and move timeouts,
`kStall`, `kHomingStall`) counts all of it, so a stall can trip them early.
Two periods (`ObservationGap` in `params.h`) are at most the owner timeout
in any config the loader accepts; a gap of exactly two periods (one missed
tick) is observed time. A hold, which drives rather than permits, keeps its latch until
`HardwareLink::output_interruptions()` advances (a gateway boot or epoch
change, such as a command expiry, or a request gap longer than the node's
owner timeout), and is taken again only then (`hold()` below).

Each class allocates only in its constructor. A bad parameter throws
`std::invalid_argument` naming `<name>.<key>` at construction. By then the
constructor has opened its devices (the motor, so the node's hardware
request and flush; `PositionMechanism` a Driver Station reader), which stay
on the node. From Python (`talos.mechanisms`) the error raises `TalosError`
with that message, and the node then never starts, even if it caught the
error: its start (`sim.add`, `talos.run`, `--describe`) fails naming the
class and the error, as for a
[hosted class](../../docs/NODE_DEVELOPMENT_GUIDE.md#c-nodes-hosted-from-python).

## PositionMechanism

Positions are mechanism rotations as the motor reports them, in its position
frame (NODE_DEVELOPMENT_GUIDE.md "Rezero and position frames"). Phases:
`kUnhomed`, `kHoming`, `kReady`, `kMoving`, `kAtGoal`, `kFaulted`.
`state()` is `control::PositionState`: `goal_rot` is 0 whenever no goal is
driven, and `enabled` (`driving()`) is false whenever nothing is driven, so
a homing push is `enabled` with `goal_rot` 0.

`at_goal()` (`kAtGoal`) says the mechanism is within `tolerance_rot` of
this tick's `goal_rot()`, not of what the consumer asked for, on a recent
position sample at this tick (`Motor::position_age()` plus
`HardwareLink::age()` at most `ReadinessAgeBound`, four status periods, 20 ms
at 200 Hz; an unknown or older sample drops `at_goal()` and restarts
`at_goal_debounce_us` while continuing to drive, REQ-DEV-22). Under
`hold()` that goal is the latch, so a hold is at goal where it began, and
after a re-latch (below) at the sagged position: with the default
`at_goal_debounce_us = 0` that is the first tick back. A consumer that acts
on reaching a particular position also compares `goal_rot()` with it, as
the example superstructure's `elevator_at` does
([examples/superstructure](../../examples/superstructure/cpp/superstructure.h)).

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `tolerance_rot` | rot | required, > 0 | at goal within this |
| `at_goal_debounce_us` | µs | 0 | continuously in tolerance this long before `kAtGoal`, counting at most two node periods between ticks; leaving is immediate |
| `min_rot`, `max_rot` | rot | -inf, +inf | goals clamp to this travel (after wrap); required and finite when `wrap_rot > 0` or `homing` is not `"none"` |
| `units_per_rot` | your unit / rot | 1 | for `set_goal_units()` and `position_units()` |
| `wrap_rot` | rot | 0 (off) | a goal goes to its equivalent (`goal + k * wrap_rot`) nearest the current position, inside the travel when one is: a turret (whose finite travel keeps it from winding its cables) |
| `control` | | `"motion_magic"` | or `"position"` (plain position PID) |
| `slot` | | 0 | the controller gain slot, 0 to 2 |
| `gravity` | | `"elevator"` | `"elevator"`: `+gravity_v` always; `"arm"`: `gravity_v * cos(2π (position - gravity_zero_rot))` |
| `gravity_v` | V | 0 | added to the target's feedforward; refused at construction while the motor's `slot<slot>` `g` is nonzero (one gravity source) |
| `gravity_zero_rot` | rot | 0 | arm position where it is level on the positive side |
| `homing` | | `"none"` | see below |
| `stall_time_us` | µs | 0 (off) | short of the goal with `|velocity| <= stall_velocity_rps` and `|current| >= stall_current_a` this long: fault `kStall` |
| `stall_velocity_rps` | rot/s | 0.05 | |
| `stall_current_a` | A | 0 | 0 judges by velocity alone |
| `move_timeout_us` | µs | 0 (off) | continuously outside `tolerance_rot` of one goal this long: fault `kMoveTimeout` (a goal change beyond `tolerance_rot` or any tick within `tolerance_rot` restarts the timer, so holding at goal does not time out on a later perturbation, and boundary oscillation across `tolerance_rot` refreshes it) |

Homing sets the frame; until it holds the mechanism drives no goal. Only
`set_goal()` starts homing: `hold()` on an unhomed mechanism is neutral
(`kUnhomed`), since there is no position to hold. A homing `rezero` that
`Motor::rezero` refuses for a late motor position, or an absolute homing
whose two samples are too far apart (both `RezeroAgeBound`, NODE_DEVELOPMENT_GUIDE.md
"Rezero and position frames"), leaves the mechanism unhomed and is retried
on the next tick; a stall push keeps pushing meanwhile.

| `homing` | Frame from | Keys |
|---|---|---|
| `"none"` | the motor's absolute frame; construction refuses a `"rezero"`-frame motor, which would never drive | |
| `"limit_switch"` | `rezero(home_rot)` after `home_samples` consecutive closed readings while unzeroed; zeroes an idle mechanism too. A switch sample that is not `connected()` (an input not answering, a gateway configuring) is no reading: it does not count, and it ends a run of closed readings, as a disconnected motor ends a homing push. Homing then completes only once the mechanism is at rest (see settling below) | `limit_switch` (digital input name), `limit_switch_closed_reads` (bool, default false: normally open to ground behind the pull-up, so a cut wire reads open), `home_samples` (default 3), `home_margin_rot` (> 0 and less than the travel from `home_rot` to the far limit), plus the drive keys |
| `"stall"` | `rezero(home_rot)` once the push has held the mechanism still (`|velocity| < homing_stall_rps`) under load (`|current()| >= homing_stall_current_a`, stator amps) for `homing_stall_us` (counting at most two node periods per tick), counted only once the current push has moved it `homing_min_travel_rot` in `homing_v`'s direction (toward `home_rot`) from where that push began or has lasted `homing_min_push_us`, so a slow start is not taken for the stop; a goal lost mid-push ends the push, and its motion does not count for the next; so does an advance of `HardwareLink::output_interruptions()` (a gateway neutral or a request gap past the node's owner timeout), while tick jitter within the owner timeout keeps the powered push running so stall homing still succeeds; and a one-tick position step faster than the motor's `max_velocity_rps` allows (a frame jump, not motion) starts the push over | the drive keys, `homing_stall_current_a` (A, required, > 0 and below the motor's `stator_limit_a`), `homing_min_push_us` (µs, required, > 0), `homing_min_travel_rot` (rot, required, > 0 and less than the travel); `homing_timeout_us` must exceed `homing_min_push_us + homing_stall_us` plus two node periods. Since stillness under load after the minimum push is taken as the stop, `homing_v` must be enough to move the mechanism against its worst-case load (friction, gravity, a held piece) anywhere in its travel; a push too weak to move it homes wherever it sticks |
| `"absolute"` | `rezero(sensor * absolute_rot_per_sensor_rot + absolute_offset_rot)` whenever unzeroed and both read, with sample ages at the same State (`position_age()`) known and at most `RezeroAgeBound` apart (so without waiting for the bridge's clock mapping), without motion | `absolute_sensor` (CANcoder name), `absolute_rot_per_sensor_rot` (default 1), `absolute_offset_rot` (rot, default 0), `absolute_margin_rot` (rot, required, > 0). The RoboRIO configures every CANcoder's discontinuity at 0.5, so it reads absolute position in [-0.5, 0.5) rotations (`PhoenixBackend.cpp`); the frame can name only the one sensor rotation `absolute_offset_rot ± 0.5·|absolute_rot_per_sensor_rot|`. The whole physical range must lie strictly inside it: the travel `min_rot..max_rot` widened by `absolute_margin_rot` at each end, which must cover the hard stops and any overshoot past the travel, since a mechanism resting just past the window reads across the discontinuity and takes a frame a whole sensor rotation away. `SimHardware` and the physics simulator wrap a CANcoder reading the same way |

Stall homing reads stator current. Component tests set it with
`SimHardware::set_motor(..., stator_current_a)`. The physics simulator
(`sim_gateway --physics`) models it as a winding, (applied volts - back-EMF)
over the motor's resistance, clamped to `stator_limit_a` (fed back into rotor
dynamics), so it peaks at stall and falls with speed: a 1 V homing push into
a `[[simulation.hard_stops]]` stop draws about 30 A on a Kraken X60, and stall
homing with a realistic `homing_stall_current_a` homes there
(`stall_homing_sim_test`). Limit-switch homing homes against the physics backend's home
switch (`PhysicsSimBackend::SetHomeSwitches`, talOS/hardware/README.md
"Simulation Backends"), which closes at a configured position of the motor.

The switch sets the frame wherever the mechanism is when the run of closed
readings completes, usually still moving at the homing speed, and the switch
need not be at a hard stop. A profiled move started then would begin at that
speed and overshoot past the switch by about v² / (2 × `acceleration_rps2`).
So a limit-switch mechanism settles first: it stays unhomed (`homed()` false;
`kHoming` with `driving()` false on a live goal, `kUnhomed` otherwise),
commanding neutral (the motor's `brake` or coast), until its last
`home_samples` velocity samples with valid feedback were all slower than
`homing_stall_rps`; an invalid reading breaks the run, and so does a late
one, whose velocity was more than `RezeroAgeBound` (two status periods, 10 ms
at 200 Hz) old at its State (`Motor::velocity_age()`): during a CAN gap the
gateway repeats the last velocity, valid until `command_timeout_us`, and one
slow sample must not count as rest on every tick of the gap. A sample counts
once however many ticks read it (a node faster than the gateway reads each
State twice; a repeated sample is still recent for two status periods): it is
new when its acquisition time (its State's publication less its age) is more
than half a status period after the last one's, and a new sample taken for a
repeat only delays homing. New samples count on any tick, enabled or not,
with or without a goal, and before the zero too, so a mechanism already at rest when the switch zeroes it (against a stop, or
resting on its switch at power-on) is homed at once. On a live goal the
settling is bounded by `homing_timeout_us`, counted from its first live tick
after the zero: one that
never comes to rest (back-driven, falling) faults `kHomingTimeout`. A Driver
Station disable while settling ends the homing run as during the push: the
timeout starts over. Stall homing sets its frame only on stillness, and
absolute homing does not move the mechanism, so neither settles.

Drive keys, all required except `home_rot`: `homing_v` (V, nonzero, at most
half the motor's `max_voltage`, pointing at `home_rot`, which must be the
travel end that way: `min_rot` for a negative `homing_v`, `max_rot` for a
positive one), `home_rot` (rot, default 0), `homing_timeout_us` (> 0),
`homing_stall_rps` (rot/s, > 0), `homing_stall_us` (> 0). Homing drives
`homing_v` only on a live goal; losing the goal ends the push (its motion
evidence starts over with the next) but not the timeout, which counts from the first push since the last zero or Driver
Station disable (for settling, since the zero or a disable). The timeout always faults; it never homes. A device reset or
a RoboRIO reboot that drops the zero sends the mechanism back to homing.

Faults latch neutral (`kFaulted`) until `clear_fault()` or a Driver Station
that reports disabled; a stale link does not clear them:
`kHomingTimeout`; `kHomingStall` (limit-switch homing pushed a mechanism
slower than `homing_stall_rps` for `homing_stall_us`); `kSwitchStuck` (the
switch reads closed, on a valid sample, with the homed mechanism more than
`home_margin_rot` into its travel); `kStall`; `kMoveTimeout`.

`hold()` drives to the position the mechanism had when the current run of
`hold()` calls began; it too needs a live target. When
`HardwareLink::output_interruptions()` advances (a gateway boot or epoch
change such as a command expiry, or a request gap longer than the node's
owner timeout), outputs may have gone neutral and the mechanism may have
sagged unseen: if it now reads more than `tolerance_rot` from the latch,
`hold()` re-latches where it is rather than driving it back; within
tolerance it keeps the latch. Without an output interruption the latch
stands however far the mechanism reads from it, so a node ticking
persistently past two periods within its owner timeout does not walk the
latch down by the hold's steady-state error.

A node whose ticks land persistently more than its owner timeout apart is
sent neutral by the bridge in every gap (advancing `output_interruptions()`
each tick), so whenever the mechanism reads
more than `tolerance_rot` from the latch on the tick back (the hold's
steady-state error plus what it sagged) the hold is taken again where it
reads (clamped to the travel), every tick: the latch walks by that error
each tick, the way the mechanism sags, until `min_rot` or `max_rot` or a
stop, while `/hw/status` raises `alert_warning_owner_timed_out`.

## Writing the arm yourself

A node may drive its `Motor` directly instead. Then the cases the library
handles for you are yours: owning the node means owning them. An arm that
homes on a switch must at least bound its push toward the switch, check
that the switch opens when the arm leaves it, latch a failure, and push
gently. To start from a node that does all four in your own code, scaffold
the arm with `--raw`, from a robot repository:

```sh
bazel run @talos//tools:new_subsystem -- arm --lang cpp --type position --raw
```

Every line of the homing and limits is then in `arm/arm.h` (`arm.py` with
`--lang py`, line for line the same), on the node's own `Motor`, home
switch `arm_home` and `talos::DriverStation`; the package does not depend
on `talOS/mechanisms`. The summary line adds `Written with --raw: every
line of homing and limits written in your own file, with its tests.`

The node zeroes the motor on the switch once the arm is at rest
(`Motor::rezero`), then runs Motion Magic to the goal inside a fixed
travel, and reports `FAILED` in `ArmState`'s `homing` field on either fault
below. It reads the Driver Station only to clear a failure. The constants at
the end of the class (`kMaxRot`, `kHomingVolts`, `kMaxPushTicks`,
`kHomeMarginRot`; upper case at the top of the Python file) are
placeholders sized for the simulation; set each for your mechanism:

- **The push is bounded.** A switch that never closes (a cut wire reads
  open) would otherwise push the arm into its bottom stop for as long as
  the button is held. In the simulation the push moves the arm about
  4 rot/s, so it crosses the 2-rotation travel (`kMaxRot`) and the 0.1
  rotations to the switch in about half a second; `kMaxPushTicks` allows
  twice that. On your mechanism, time a push across the full travel at
  `kHomingVolts` and allow about twice that, in ticks of the subsystem's
  `period_us`. The bound counts every push since the last zero or
  disable: releasing the button and pressing again does not start a new
  one.
- **A stuck switch is caught early.** A switch stuck or shorted closed
  with the arm mid-travel at power-on zeroes the arm there, and Motion
  Magic would then take it up to `kMaxRot` past the real top. So after
  each zero, the arm goes no farther than `kHomeMarginRot` above it until
  the switch has read open; still closed within 0.05 of that, the switch
  cannot be right, and the arm fails. That is what is not caught: from a
  wrong zero the arm can still move up to `kHomeMarginRot`, which from a
  zero near the top is into the far stop, at the stator limit. Keep
  `kHomeMarginRot` as small as your switch allows: the distance from
  the zero at which it reliably opens, plus a little. In the simulation
  it opens about 0.06 rotations up.
- **Failed stays failed** (neutral) until the Driver Station reports
  disabled. Releasing the button, a stale lane, a non-finite target or a
  motor that briefly reads disconnected does not clear it, so none of
  them starts another push into the stop. `Target::get()` returns null for
  a release and a stale lane alike, so the node cannot tell them apart.
- **The push is gentle.** `kHomingVolts` is low, and the motor's
  `stator_limit_a` bounds how hard any command, the push included, can
  drive the arm into a stop. The subsystem file sets a provisional 20 A,
  not the motor's 80 A; choose the real value for your mechanism. Soft
  limits do not bound this travel: they stay in the motor's power-on
  frame, which a rezero does not move, and config load refuses them
  unless `position_frame = "absolute"`.

The subsystem file has no `[arm]` table, and the `Next:` simulation block
no `[subsystems.arm.arm]`: those keys are the library's parameters, and
the launcher refuses a key no node reads. `node_test.cc` carries the node
test matrix, with goals inside the travel, and six tests of the node's
own homing and limits: `HomingThatNeverReachesTheSwitchFails`,
`FailureLatchesUntilDisabled`, `ShortPressesShareOnePushBound` (five
0.3 s presses push for at most `kMaxPushTicks` in all),
`StuckSwitchStopsWithinTheMargin`,
`GoalOutsideTheTravelClampsToIt` (goals of 5.0 and -1.0 demand 2.0 and 0)
and `ZeroWaitsForRest` (no zero while the motor still moves on the
switch). The
fixture starts the arm on its switch (closed); `StartOffHome()` opens it.
`hw.ideal_motors()` makes the simulated motor reach each demand at once,
so in `StuckSwitchStopsWithinTheMargin` the switch, never opened, is still
closed with the arm 0.15 above a zero taken 1.9 rotations up its travel. The tests' times and
positions follow the constants: change them together. The
[mechanisms README](#positionmechanism)
treats each case more fully (homing stall checks, settling, timeouts).

Its `Next:` prints a simulation block for `robot_sim.toml` and the
launcher command that runs it with the arm's button held. To see the
bounded push, set `sim_closed_at_rot = -10.0` in that block, a switch the
push never reaches, run that command, and read the session it prints
([first mechanism](../../docs/FIRST_MECHANISM.md#4-make-it-move-in-simulation)
has the walk; here the arm held button 6, `buttons=32`):

```sh
bazel run @talos//talOS/launcher:log_dump -- --node arm --topic /arm/state /tmp/talos_logs/<session> \
  | grep -E 'enabled: true|FAILED' | awk 'NR%10==1' | head -7
```

```text
      arm.ArmState {enabled: true, position_rot: 0, connected: true, at_goal: false, homing: HOMING}
      arm.ArmState {enabled: true, position_rot: -0.6280817140569875, connected: true, at_goal: false, homing: HOMING}
      arm.ArmState {enabled: true, position_rot: -1.4583854001985153, connected: true, at_goal: false, homing: HOMING}
      arm.ArmState {enabled: true, position_rot: -2.29171139162933, connected: true, at_goal: false, homing: HOMING}
      arm.ArmState {enabled: true, position_rot: -3.12503989562298, connected: true, at_goal: false, homing: HOMING}
      arm.ArmState {enabled: false, position_rot: -3.9583273858280004, connected: true, at_goal: false, homing: FAILED}
      arm.ArmState {enabled: false, position_rot: -4.041465745773393, connected: true, at_goal: false, homing: FAILED}
```

It pushed for one second, stopped and reported `FAILED`, neutral, and still
reported `FAILED` after the button was released: only a disable clears it.
Put `sim_closed_at_rot` back to `-0.1` afterwards.

## VelocityMechanism

Velocities are mechanism rot/s. Goals clamp to the motor's own
`max_velocity_rps`. Phases: `kStopped`, `kSpinningUp`, `kAtSpeed`. `state()`
is `control::VelocityState` (`requested_rps` is the clamped goal).

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `at_speed_entry_rps` | rot/s | 2.0 | entry band around the clamped goal |
| `at_speed_entry_tick_count` | ticks | 3 | consecutive ticks in the entry band, none after a node stall but the first, to become at speed |
| `at_speed_exit_frac` | fraction | 0.1, in (0, 1] | stays at speed while the error is within `max(at_speed_entry_rps, at_speed_exit_frac * |goal|)` |
| `spin_down_rps2` | rot/s² | 0 (off) | a live goal smaller than (or opposite to) the last command is approached at most this fast; losing the goal is neutral at once, and the first goal after a tick that drove nothing (a lost goal, a disable, a node start, more than two node periods since the last driving tick, or an advance of `HardwareLink::output_interruptions()`, i.e. a gateway neutral or owner timeout) is approached from the measured velocity, so a wheel that kept spinning is not reversed at once, nor a braking one spun back up toward an old command. Two periods are at most the owner timeout in any config the loader accepts (an actuator owner's `period_us` is at most a quarter of `command_timeout_us`, so the owner timeout is half of it); a gap of exactly two periods (one missed tick) without an output interruption continues the ramp, and a tick restarting after a longer gap or output interruption steps one node period at this rate toward the goal from the measured velocity, so a node whose ticks land persistently past two periods (an overrunning `update()`) still winds the wheel down, and a long stall gives no jump. Only from a finite sample at most `ReadinessAgeBound` old at that tick (`Motor::velocity_age()` plus `HardwareLink::age()`), since a frame frozen by a CAN gap, or a State by a link gap, stays valid while a braking wheel slows; without one the tick drives nothing (neutral, `kStopped`) and the next tries again, so the first goal waits for a recent sample; construction refuses `spin_down_rps2 > 0` when `[robot] period_us >= ReadinessAgeBound`, naming `<name>.spin_down_rps2`, rather than silently holding the first goal neutral |
| `slot` | | 0 | gain slot |

A goal of at most 1e-3 rot/s is never at speed, and a change of the clamped
goal by more than 1e-3 rot/s restarts the entry count (asked goals beyond
`max_velocity_rps` that clamp to the same goal do not). So does a driving
tick more than two node periods after the last (a stalled node), or an
advance of `HardwareLink::output_interruptions()` (a gateway neutral or
owner timeout): it loses
at speed and counts as the first entry tick, so a node ticking persistently
that far apart is at speed only with an `at_speed_entry_tick_count` of 1,
even with the wheel at speed and its demand kept by the bridge (a gap
within the owner timeout): at speed is a permit, and the time between such
ticks was not observed. A tick counts
toward at speed only on a recent velocity sample at this tick:
`Motor::velocity_age()` plus `HardwareLink::age()` at most `ReadinessAgeBound`
(`devices.h`: four status periods,
20 ms at 200 Hz, the age at which the RoboRIO reports a signal late; wider
than `RezeroAgeBound` so one late frame does not flap readiness). That sum uses
the State's sample age and the node's own clock, so at speed does not wait for
the bridge's clock mapping. Any other sample, an unknown age included, loses at
speed and restarts the entry count.
During a CAN or link gap the gateway or link keeps reporting the last velocity,
valid until its age reaches `command_timeout_us`; this rule keeps a frozen
in-band reading from holding at speed. The 2026 robot's shooter (in that robot's
repository) is one `VelocityMechanism`, keyed by its `[flywheel]` table.
`VelocityMechanism` drives nothing with a disconnected motor.

## RollerWithSensor

A voltage roller and a digital piece sensor. Commands: `kIdle`, `kIntake`,
`kEject`, `kFeed`. Phases: `kIdle` (neutral), `kIntaking` (`intake_v` until
a piece), `kHolding` (`hold_v`, or neutral without one, while the piece
stays), `kEjecting` (`eject_v` for `eject_us`), `kFeeding` (`feed_v` for
`feed_us`). A run starts from `kIntaking` or `kHolding` when asked, and from
`kIdle` only with `idle_runs` and only when newly asked: a command that
differs from the last tick's request, where a tick with no live request (a
release or a stale lane) counts as `kIdle`. A held button runs once; press,
release, press runs twice. Refusing a press held through a disable or a
stale spell is the producer's job (`talos::OperatorArming`, which teleop
producers use). With no
live request the roller is neutral and the phases carry on as if asked for
`kIdle`: a held piece stays `kHolding` and a timed run finishes its clock.
Losing enable (`robot_enabled` false: a Driver Station disable, a stale
link) cancels intaking and any timed run, back to `kIdle`, so a re-enable
within `eject_us` does not resume it; a held piece stays `kHolding`.

A piece sensor sample that is not `connected()` (an input not answering, a
gateway configuring, a stale link) is no reading, whatever value it carries:
`has_piece()` keeps its last valid value (false before the first), and a run
of piece readings still inside `sensor_debounce_us` starts over, so only
consecutive valid readings complete the debounce. While it lasts
`sensor_connected()` is false and `kIntaking` is neutral (it stops on the
sensor, and a piece may arrive meanwhile); `kHolding` keeps `hold_v` on the
piece it last saw, and a timed `kEjecting` or `kFeeding` runs on, since
neither needs the sensor to stop. An owner can publish `sensor_connected()`
beside the phase.

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `sensor` | | required | the `[digital_inputs]` name |
| `sensor_inverted` | | false | true when the input reads false with a piece |
| `sensor_debounce_us` | µs | 0 | a piece must read this long before `has_piece()`, counting at most two node periods between readings; losing it is immediate |
| `intake_v` | V | required | |
| `hold_v` | V | none (neutral) | |
| `eject_v` | V | required | |
| `eject_us` | µs | required, > 0 | |
| `feed_v` | V | `intake_v` | |
| `feed_us` | µs | `eject_us` | |
| `idle_runs` | | false | an eject or feed newly asked in `kIdle` starts a run |

The roller reads no motor feedback: a motor whose feedback is invalid is
neutralized by the gateway, not by the roller.

## Tests

```sh
bazel test //talOS/mechanisms:all
```

One component test per class under `testing::Sim` and `SimHardware`, with
the library's share of the node test matrix (docs/TESTING.md §7), requests
refused outside `update()` and dropped after a skipped one, and each
feature: stall homing (a stop after motion, never moving, a slow start, the
timeout, succeeding across >2-period tick jitter within owner timeout while
resetting on `output_interruptions()` / gateway neutral), absolute homing (including a reset, before the clock mapping
converges, and refusing misaligned or unknown ages), upward limit-switch homing and
a stuck switch, an invalid switch sample (neither homing nor stuck), homing
paused without a goal, hold on an unhomed mechanism, stall and limit-switch
homing on the physics simulator's motor and home switch, settling after
limit-switch homing (no overshoot past a switch with no hard stop on the
physics simulator, a timeout when it never comes to rest, a disable ending
the run), gravity for elevator and arm, a hold after a node stall or gateway neutral (re-latched on `HardwareLink::output_interruptions()`, including a gateway command expiry during a short gap or caused by another owner, kept through persistent gaps within the owner timeout, and walking by its error under persistent gaps past it), turret wrap, at-goal and at-speed edges (the at-goal debounce, at speed across a node stall or gateway neutral without a tick gap, and never at speed under persistent gaps with an entry count above 1)
(including `at_goal` and `at_speed` lost when sample age plus `HardwareLink::age()`
exceeds `ReadinessAgeBound` or sample age is unknown, and reached before the
clock mapping converges, REQ-DEV-22), spin-down (including a first goal held neutral until its sample is recent at the tick, and a ramp restarted one step from the wheel after a node stall, or on every tick of a node whose ticks land persistently past two periods), faults, the roller's phases, an invalid piece-sensor sample
(a held piece kept, intaking neutral, a debounce started over), the piece
debounce across a node stall, a disable
cancelling a timed run, and a held eject running once while release-then-press runs again. Downward limit-switch homing and the
travel clamp are also tested through `examples/superstructure`'s elevator.
The tests carry the tags of REQ-SAFE-36 (`PositionMechanism`), REQ-SAFE-37 (`VelocityMechanism`) and
REQ-SAFE-38 (`RollerWithSensor`). `//talOS/python:mechanisms_test` proves
only that `talos.mechanisms` reaches these classes (requests, state, errors,
a stale lane and a disable); the behaviour is proven here once.
